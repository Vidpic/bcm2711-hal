//! The host controller: register access, clocking, resets and command issue.

use super::regs::*;
use super::{BusWidth, CardInfo, Config, Error, SdhciInstance};
use crate::arch_timer::{self, Duration, Instant};
use crate::mailbox::{self, Clock};
use crate::pac::Mmio;
use fugit::HertzU32;

// --- The host ----------------------------------------------------------------

/// An SDHCI host with (after [`Sdhci::init_card`]) a card.
#[derive(Debug)]
pub struct Sdhci<I: SdhciInstance> {
    pub(super) instance: I,
    pub(super) regs: Mmio,
    pub(super) config: Config,
    pub(super) base_hz: u32,
    pub(super) clock_hz: u32,
    pub(super) v3: bool,
    pub(super) caps: u32,
    pub(super) last_write: Instant,
    pub(super) card: Option<CardInfo>,
}

impl<I: SdhciInstance> Sdhci<I> {
    /// Resets the controller, powers the slot at 3.3 V and sets the
    /// identification clock. Does not talk to the card yet.
    pub fn new(instance: I, config: Config) -> Result<Self, Error> {
        let regs = I::regs();
        let version = (regs.read(SLOT_VERSION) >> 16) & 0xFF;
        let caps = regs.read(CAPABILITIES);
        let base_hz = match config.base_clock {
            Some(hz) => hz.raw(),
            None => firmware_clock(I::CLOCK).unwrap_or(((caps >> 8) & 0xFF) * 1_000_000),
        };
        if base_hz == 0 {
            return Err(Error::NoBaseClock);
        }
        let mut host = Self {
            instance,
            regs,
            config,
            base_hz,
            clock_hz: 0,
            v3: version >= 2,
            caps,
            last_write: arch_timer::now(),
            card: None,
        };
        host.reset_host()?;
        Ok(host)
    }

    /// Releases the controller.
    pub fn free(self) -> I {
        self.instance
    }

    /// Base clock of the controller in Hz.
    pub fn base_clock(&self) -> HertzU32 {
        HertzU32::from_raw(self.base_hz)
    }

    /// SDHCI specification version field (0 = 1.00, 1 = 2.00, 2 = 3.00).
    pub fn spec_version(&self) -> u8 {
        ((self.regs.read(SLOT_VERSION) >> 16) & 0xFF) as u8
    }

    /// Card-detect bit (unreliable on boards with `broken-cd`).
    pub fn card_present(&self) -> bool {
        self.regs.read(PRESENT_STATE) & PS_CARD_INSERTED != 0
    }

    /// Whether the write-protect switch (SD cards only) allows writing.
    pub fn write_enabled(&self) -> bool {
        self.regs.read(PRESENT_STATE) & PS_WRITE_ENABLED != 0
    }

    /// The initialised card, if any.
    pub fn card(&self) -> Option<&CardInfo> {
        self.card.as_ref()
    }

    /// Capacity of the initialised card in blocks (0 without card).
    pub fn num_blocks(&self) -> u64 {
        self.card.map_or(0, |c| c.num_blocks)
    }

    // --- register access ---

    /// Waits out the write spacing the Arasan needs (see module docs).
    fn write_spacing(&self) {
        let ns: u64 = if self.clock_hz == 0 || self.clock_hz <= 400_000 {
            6_000
        } else {
            (2_000_000_000u64 / self.clock_hz as u64).max(1_000)
        };
        let gap = Duration::from_ticks(ns * arch_timer::FREQUENCY_HZ as u64 / 1_000_000_000 + 1);
        arch_timer::wait_until(self.last_write + gap);
    }

    fn write(&mut self, offset: usize, value: u32) {
        self.write_spacing();
        self.regs.write(offset, value);
        self.last_write = arch_timer::now();
    }

    fn read(&self, offset: usize) -> u32 {
        self.regs.read(offset)
    }

    /// Read-modify-write of `mask` bits in the word holding `reg`. The reset
    /// byte of 0x2C is never written back (it self-clears).
    fn modify(&mut self, reg: usize, mask: u32, value: u32) {
        let (word, shift) = word_of(reg);
        let mut old = self.read(word);
        if word == CLOCK_WORD {
            old &= 0x00FF_FFFF;
        }
        let new = (old & !(mask << shift)) | ((value & mask) << shift);
        self.write(word, new);
    }

    fn wait_for(&self, timeout: Duration, mut done: impl FnMut(u32) -> bool, reg: usize) -> bool {
        let start = arch_timer::now();
        loop {
            if done(self.read(reg)) {
                return true;
            }
            if arch_timer::now() - start > timeout {
                return false;
            }
        }
    }

    // --- controller control ---

    pub(super) fn reset_host(&mut self) -> Result<(), Error> {
        self.software_reset(RESET_ALL)?;
        self.write(INT_ENABLE, INT_ENABLE_ALL);
        self.write(INT_SIGNAL, 0);
        self.write(INT_STATUS, 0xFFFF_FFFF);
        // 1-bit, normal speed; then 3.3 V, then bus power: the voltage must
        // be selected before SD Bus Power is set (SD Host Controller spec
        // 3.00, 2.2.11 Power Control Register; Linux sdhci_set_power does
        // the same two writes). 2 ms for the supply to settle, as Circle
        // waits on the Pi 4.
        self.modify(HOST_CTRL_WORD, 0xFFFF, POWER_330);
        self.modify(HOST_CTRL_WORD, 0xFFFF, POWER_330 | POWER_ON);
        arch_timer::wait(Duration::millis(2));
        self.modify(CLOCK_WORD + 2, 0xFF, TIMEOUT_MAX >> 16);
        self.set_clock(400_000.max(I::MIN_CLOCK_HZ))?;
        Ok(())
    }

    fn software_reset(&mut self, which: u32) -> Result<(), Error> {
        let (word, _) = word_of(CLOCK_WORD + 3);
        let keep = self.read(word) & 0x00FF_FFFF;
        self.write(word, keep | which);
        if self.wait_for(Duration::millis(100), |v| v & which == 0, word) {
            Ok(())
        } else {
            Err(Error::ResetTimeout)
        }
    }

    /// Sets the SD clock to at most `hz` and returns the rate set.
    pub(super) fn set_clock(&mut self, hz: u32) -> Result<u32, Error> {
        let hz = hz.max(I::MIN_CLOCK_HZ);
        let (field, actual) = clock_divider(self.base_hz, hz, self.v3);
        // SD clock off, new divider with the internal clock on.
        self.modify(CLOCK_WORD, 0xFFFF, 0);
        self.modify(CLOCK_WORD, 0xFFFF, field | CLK_INT_EN);
        if !self.wait_for(
            Duration::millis(20),
            |v| v & CLK_INT_STABLE != 0,
            CLOCK_WORD,
        ) {
            return Err(Error::ClockTimeout);
        }
        self.modify(CLOCK_WORD, 0xFFFF, field | CLK_INT_EN | CLK_SD_EN);
        self.clock_hz = actual;
        Ok(actual)
    }

    pub(super) fn set_bus_width(&mut self, width: BusWidth) {
        let bits = match width {
            BusWidth::One => 0,
            BusWidth::Four => HC_4BIT,
            BusWidth::Eight => HC_8BIT,
        };
        self.modify(HOST_CTRL_WORD, HC_4BIT | HC_8BIT, bits);
    }

    pub(super) fn set_high_speed(&mut self) {
        if !I::ARASAN {
            self.modify(HOST_CTRL_WORD, HC_HIGH_SPEED, HC_HIGH_SPEED);
        }
    }

    // --- commands ---

    fn decode_error(status: u32, cmd: u8) -> Error {
        let e = status >> 16;
        if e & (1 << 0) != 0 {
            Error::CommandTimeout(cmd)
        } else if e & (1 << 1) != 0 {
            Error::CommandCrc(cmd)
        } else if e & (1 << 2) != 0 {
            Error::CommandEndBit(cmd)
        } else if e & (1 << 3) != 0 {
            Error::CommandIndex(cmd)
        } else if e & (1 << 4) != 0 {
            Error::DataTimeout
        } else if e & (1 << 5) != 0 {
            Error::DataCrc
        } else if e & (1 << 6) != 0 {
            Error::DataEndBit
        } else if e & (1 << 7) != 0 {
            Error::CurrentLimit
        } else if e & (1 << 8) != 0 {
            Error::AutoCmd12
        } else {
            Error::Controller(status)
        }
    }

    /// Resets the CMD and DAT lines after an error.
    fn recover(&mut self) {
        let _ = self.software_reset(RESET_CMD | RESET_DATA);
        self.write(INT_STATUS, 0xFFFF_FFFF);
    }

    /// Issues `index` with `arg`; for data commands sets up the transfer
    /// (the caller then moves the data). Returns the response registers.
    pub(super) fn command(
        &mut self,
        index: u8,
        arg: u32,
        resp: Resp,
        data: Option<DataSetup>,
    ) -> Result<[u32; 4], Error> {
        let mut inhibit = PS_CMD_INHIBIT;
        if data.is_some() || resp == Resp::R1b {
            inhibit |= PS_DAT_INHIBIT;
        }
        if !self.wait_for(Duration::millis(500), |v| v & inhibit == 0, PRESENT_STATE) {
            self.recover();
            return Err(Error::Busy);
        }
        self.write(INT_STATUS, 0xFFFF_FFFF);

        let mut mode = 0;
        let mut flags = resp.flags() | (index as u32) << 8;
        if let Some(d) = data {
            flags |= CMD_DATA;
            mode = TM_BLOCK_COUNT_EN;
            if d.blocks > 1 {
                mode |= TM_MULTI | TM_AUTO_CMD12;
            }
            if d.read {
                mode |= TM_READ;
            }
            self.write(BLKSIZECNT, d.blocks << 16 | d.block_size);
        }
        self.write(ARGUMENT, arg);
        // Transfer mode and command in one 32-bit write (see module docs).
        self.write(CMDTM, flags << 16 | mode);

        let ok = self.wait_for(
            Duration::millis(500),
            |s| s & (INT_CMD_DONE | INT_ANY_ERROR) != 0,
            INT_STATUS,
        );
        let status = self.read(INT_STATUS);
        if !ok {
            self.recover();
            return Err(Error::Timeout);
        }
        if status & INT_ANY_ERROR != 0 {
            self.recover();
            return Err(Self::decode_error(status, index));
        }
        self.write(INT_STATUS, INT_CMD_DONE);
        let r = [
            self.read(RESP0),
            self.read(RESP0 + 4),
            self.read(RESP0 + 8),
            self.read(RESP0 + 12),
        ];

        if resp == Resp::R1b && data.is_none() {
            // Busy end: TRANSFER_COMPLETE, or DAT0 released (BROKEN_R1B).
            let ok = self.wait_for(
                Duration::millis(2000),
                |_| {
                    let s = self.regs.read(INT_STATUS);
                    let p = self.regs.read(PRESENT_STATE);
                    s & (INT_XFER_DONE | INT_ANY_ERROR) != 0
                        || (p & PS_DAT_ACTIVE == 0 && p & PS_DAT0_LEVEL != 0)
                },
                INT_STATUS,
            );
            let status = self.read(INT_STATUS);
            if status & INT_ANY_ERROR != 0 {
                self.recover();
                return Err(Self::decode_error(status, index));
            }
            if !ok {
                self.recover();
                return Err(Error::Timeout);
            }
            self.write(INT_STATUS, INT_XFER_DONE);
        }
        if I::ARASAN {
            arch_timer::wait(Duration::millis(1));
        }
        Ok(r)
    }

    pub(super) fn app_command(
        &mut self,
        index: u8,
        arg: u32,
        resp: Resp,
        data: Option<DataSetup>,
    ) -> Result<[u32; 4], Error> {
        let rca = self.card.map_or(0, |c| c.rca) as u32;
        self.command(55, rca << 16, Resp::R1, None)?;
        self.command(index, arg, resp, data)
    }

    /// Waits for the interrupt bit `bit` (or an error) of a data phase.
    fn wait_data(&mut self, bit: u32, cmd: u8) -> Result<(), Error> {
        let ok = self.wait_for(
            Duration::millis(1000),
            |s| s & (bit | INT_ANY_ERROR) != 0,
            INT_STATUS,
        );
        let status = self.read(INT_STATUS);
        if status & INT_ANY_ERROR != 0 {
            self.recover();
            return Err(Self::decode_error(status, cmd));
        }
        if !ok {
            self.recover();
            return Err(Error::Timeout);
        }
        self.write(INT_STATUS, bit);
        Ok(())
    }

    /// Reads `blocks` blocks of `size` bytes from the data port into `sink`.
    pub(super) fn read_pio(
        &mut self,
        cmd: u8,
        size: usize,
        blocks: usize,
        mut sink: impl FnMut(usize, &[u8]),
    ) -> Result<(), Error> {
        let mut buf = [0u8; BLOCK_LEN];
        for i in 0..blocks {
            self.wait_data(INT_READ_READY, cmd)?;
            for chunk in buf[..size].as_chunks_mut::<4>().0 {
                chunk.copy_from_slice(&self.regs.read(DATA).to_le_bytes());
            }
            sink(i, &buf[..size]);
        }
        self.wait_data(INT_XFER_DONE, cmd)
    }

    /// Writes `blocks` blocks from `source` through the data port.
    pub(super) fn write_pio(
        &mut self,
        cmd: u8,
        blocks: usize,
        mut source: impl FnMut(usize, &mut [u8; BLOCK_LEN]),
    ) -> Result<(), Error> {
        let mut buf = [0u8; BLOCK_LEN];
        for i in 0..blocks {
            source(i, &mut buf);
            self.wait_data(INT_WRITE_READY, cmd)?;
            for chunk in buf.as_chunks::<4>().0 {
                // The data port is exempt from the write spacing.
                self.regs.write(
                    DATA,
                    u32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]),
                );
            }
        }
        self.wait_data(INT_XFER_DONE, cmd)
    }

    /// CMD13: card status.
    pub(super) fn card_status(&mut self) -> Result<u32, Error> {
        let rca = self.card.map_or(0, |c| c.rca) as u32;
        Ok(self.command(13, rca << 16, Resp::R1, None)?[0])
    }

    /// Waits until the card is back in the transfer state and ready.
    pub(super) fn wait_ready(&mut self) -> Result<(), Error> {
        let start = arch_timer::now();
        loop {
            let s = self.card_status()?;
            if s & R1_ERRORS != 0 {
                return Err(Error::CardStatus(s));
            }
            if s & R1_READY_FOR_DATA != 0 && (s >> 9) & 0xF == R1_STATE_TRAN {
                return Ok(());
            }
            if arch_timer::now() - start > Duration::millis(2000) {
                return Err(Error::Timeout);
            }
        }
    }
}

/// Reads a firmware clock, switching it on first if it is off.
fn firmware_clock(clock: Clock) -> Option<u32> {
    if mailbox::clock_enabled(clock) == Ok(false) {
        let _ = mailbox::set_clock_enabled(clock, true);
    }
    match mailbox::clock_rate(clock) {
        Ok(hz) if hz != 0 => Some(hz),
        _ => None,
    }
}

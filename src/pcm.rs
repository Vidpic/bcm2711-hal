//! PCM / I2S audio interface.
//!
//! One block with a 64-word TX FIFO and RX FIFO, two channels per frame in
//! each direction. Clock and frame sync can each be master (output) or slave
//! (input). As master, the bit clock comes from [`ClockId::Pcm`] of the
//! clock manager and must run before the interface is enabled.
//!
//! ```no_run
//! # use bcm2711_hal::{clocks::*, gpio::Pins, pac::Peripherals, pcm::*};
//! # use bcm2711_hal::fugit::RateExtU32;
//! let p = Peripherals::take().unwrap();
//! let pins = Pins::new(p.GPIO);
//! let mut cm = ClockManager::new(p.CM);
//! // 48 kHz * 2 channels * 32 bit slots = 3.072 MHz bit clock.
//! cm.enable(ClockId::Pcm, ClockSource::PlldPer, 3_072.kHz(), Mash::Stage1).unwrap();
//! let pins = (
//!     pins.gpio18.into_alt0(),
//!     pins.gpio19.into_alt0(),
//!     NoPin,
//!     pins.gpio21.into_alt0(),
//! );
//! let mut pcm = Pcm::new(p.PCM, pins, PcmConfig::i2s(16, 32)).unwrap();
//! pcm.write_blocking(&[0, 0]);
//! pcm.start_tx();
//! ```
//!
//! [`ClockId::Pcm`]: crate::clocks::ClockId::Pcm

use crate::pac::{self, Mmio, PCM, Peripheral};
use crate::typelevel::Sealed;

pub use crate::typelevel::NoPin;

const CS: usize = 0x00;
const FIFO: usize = 0x04;
const MODE: usize = 0x08;
const RXC: usize = 0x0C;
const TXC: usize = 0x10;
const DREQ: usize = 0x14;
const INTEN: usize = 0x18;
const INTSTC: usize = 0x1C;

const CS_EN: u32 = 1 << 0;
/// RAM standby release. Not in the BCM2711 datasheet (bits 31:25 shown
/// reserved); Linux `bcm2835-i2s.c` sets it in startup ("Disable STBY",
/// needs at least 4 PCM clocks to take effect), as does Circle's I2S
/// driver. Without it the FIFO RAM stays in standby.
const CS_STBY: u32 = 1 << 25;
const CS_RXON: u32 = 1 << 1;
const CS_TXON: u32 = 1 << 2;
const CS_TXCLR: u32 = 1 << 3;
const CS_RXCLR: u32 = 1 << 4;
const CS_TXTHR_SHIFT: u32 = 5;
const CS_RXTHR_SHIFT: u32 = 7;
const CS_DMAEN: u32 = 1 << 9;
const CS_TXSYNC: u32 = 1 << 13;
const CS_RXSYNC: u32 = 1 << 14;
const CS_TXERR: u32 = 1 << 15;
const CS_RXERR: u32 = 1 << 16;
const CS_TXD: u32 = 1 << 19;
const CS_RXD: u32 = 1 << 20;
const CS_TXE: u32 = 1 << 21;
const CS_RXSEX: u32 = 1 << 23;
const CS_SYNC: u32 = 1 << 24;

const MODE_FSI: u32 = 1 << 20;
const MODE_FSM: u32 = 1 << 21;
const MODE_CLKI: u32 = 1 << 22;
const MODE_CLKM: u32 = 1 << 23;
const MODE_FTXP: u32 = 1 << 24;
const MODE_FRXP: u32 = 1 << 25;
const MODE_PDME: u32 = 1 << 26;
const MODE_PDMN: u32 = 1 << 27;
const MODE_CLK_DIS: u32 = 1 << 28;
/// Gray code mode control (`PCM_GRAY` in Broadcom's `pcm.h`).
const GRAY: usize = 0x20;
const GRAY_EN: u32 = 1 << 0;
const GRAY_CLR: u32 = 1 << 1;
const GRAY_FLUSH: u32 = 1 << 2;

/// DMA request line for transmit.
pub const DREQ_TX: u8 = 2;
/// DMA request line for receive.
pub const DREQ_RX: u8 = 3;

/// Polls of the SYNC bit before giving up (the PCM clock is not running).
const SYNC_POLLS: u32 = 1_000_000;

/// A pin that can be PCM_CLK.
pub trait ClkPin: Sealed {}
/// A pin that can be PCM_FS.
pub trait FsPin: Sealed {}
/// A pin that can be PCM_DIN.
pub trait DinPin: Sealed {}
/// A pin that can be PCM_DOUT.
pub trait DoutPin: Sealed {}

macro_rules! pcm_pins {
    ($Trait:ident: $($Id:ident => $F:ident),+) => {$(
        impl<P: crate::gpio::PullType> $Trait
            for crate::gpio::Pin<crate::gpio::$Id, crate::gpio::$F, P> {}
    )+};
}

pcm_pins!(ClkPin: Gpio18 => FunctionAlt0, Gpio28 => FunctionAlt2);
pcm_pins!(FsPin: Gpio19 => FunctionAlt0, Gpio29 => FunctionAlt2);
pcm_pins!(DinPin: Gpio20 => FunctionAlt0, Gpio30 => FunctionAlt2);
pcm_pins!(DoutPin: Gpio21 => FunctionAlt0, Gpio31 => FunctionAlt2);
impl DinPin for NoPin {}
impl DoutPin for NoPin {}

/// `(clk, fs, din, dout)`; `din` or `dout` may be [`NoPin`].
pub trait ValidPinout: Sealed {}
impl<C: ClkPin, F: FsPin, I: DinPin, O: DoutPin> ValidPinout for (C, F, I, O) {}

/// Position and width of one channel in the frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ChannelConfig {
    /// First bit clock of the channel, counted from the start of the frame
    /// (0-1023).
    pub position: u16,
    /// Width in bits (8-32).
    pub width: u8,
}

impl ChannelConfig {
    /// RXC/TXC half-word for this channel (CHxWEX, CHxEN, CHxPOS, CHxWID).
    const fn bits(&self) -> u32 {
        let w = self.width as u32 - 8;
        let (wex, wid) = if w >= 16 { (1, w - 16) } else { (0, w) };
        wex << 15 | 1 << 14 | (self.position as u32 & 0x3FF) << 4 | wid
    }
}

/// Interface configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PcmConfig {
    /// Drive PCM_CLK (from the PCM clock generator); otherwise it is an
    /// input.
    pub clock_master: bool,
    /// Generate PCM_FS; otherwise lock onto the incoming frame sync.
    pub frame_master: bool,
    /// Outputs change on the falling edge, inputs are sampled on the rising
    /// edge (CLKI), as I2S needs.
    pub clock_invert: bool,
    /// Invert the frame sync (frame starts with a falling edge).
    pub frame_sync_invert: bool,
    /// Frame length in bit clocks (1-1024).
    pub frame_length: u16,
    /// Frame sync length in bit clocks (master only; 0 = off).
    pub frame_sync_length: u16,
    /// Transmit channels 1 and 2.
    pub tx: [Option<ChannelConfig>; 2],
    /// Receive channels 1 and 2.
    pub rx: [Option<ChannelConfig>; 2],
    /// Pack both 16-bit TX channels into one FIFO word.
    pub tx_packed: bool,
    /// Pack both 16-bit RX channels into one FIFO word.
    pub rx_packed: bool,
    /// Sign-extend received samples to 32 bits.
    pub rx_sign_extend: bool,
}

impl PcmConfig {
    /// Standard I2S, clock and frame master: two `sample_bits` channels in
    /// `slot_bits`-wide slots (frame = 2 slots), data one clock after the
    /// LRCLK edge, left channel while LRCLK is low.
    pub const fn i2s(sample_bits: u8, slot_bits: u16) -> Self {
        let left = ChannelConfig {
            position: 1,
            width: sample_bits,
        };
        let right = ChannelConfig {
            position: slot_bits + 1,
            width: sample_bits,
        };
        Self {
            clock_master: true,
            frame_master: true,
            clock_invert: true,
            frame_sync_invert: true,
            frame_length: 2 * slot_bits,
            frame_sync_length: slot_bits,
            tx: [Some(left), Some(right)],
            rx: [Some(left), Some(right)],
            tx_packed: false,
            rx_packed: false,
            rx_sign_extend: true,
        }
    }

    /// Like [`Self::i2s`] with clock and frame sync from the codec.
    pub const fn i2s_slave(sample_bits: u8, slot_bits: u16) -> Self {
        Self {
            clock_master: false,
            frame_master: false,
            ..Self::i2s(sample_bits, slot_bits)
        }
    }

    fn validate(&self) -> Result<(), Error> {
        if self.frame_length == 0 || self.frame_length > 1024 || self.frame_sync_length > 1023 {
            return Err(Error::BadFrame);
        }
        for ch in self.tx.iter().chain(self.rx.iter()).flatten() {
            if !(8..=32).contains(&ch.width) || ch.position > 1023 {
                return Err(Error::BadChannel);
            }
        }
        Ok(())
    }

    /// The MODE register value.
    pub const fn mode_bits(&self) -> u32 {
        let mut v = ((self.frame_length as u32).saturating_sub(1) & 0x3FF) << 10
            | (self.frame_sync_length as u32 & 0x3FF);
        if !self.clock_master {
            v |= MODE_CLKM;
        }
        if !self.frame_master {
            v |= MODE_FSM;
        }
        if self.clock_invert {
            v |= MODE_CLKI;
        }
        if self.frame_sync_invert {
            v |= MODE_FSI;
        }
        if self.tx_packed {
            v |= MODE_FTXP;
        }
        if self.rx_packed {
            v |= MODE_FRXP;
        }
        v
    }

    /// The TXC or RXC register value for two channels.
    pub const fn channel_bits(channels: &[Option<ChannelConfig>; 2]) -> u32 {
        let mut v = 0;
        if let Some(c) = &channels[0] {
            v |= c.bits() << 16;
        }
        if let Some(c) = &channels[1] {
            v |= c.bits();
        }
        v
    }
}

/// Configuration and runtime errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// Frame or frame sync length out of range.
    BadFrame,
    /// A channel width is not 8-32 or its position exceeds 1023.
    BadChannel,
    /// The SYNC bit did not echo back: the PCM clock is not running.
    NoClock,
}

/// TX FIFO level at which TXW is set (and the TX interrupt fires).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TxThreshold {
    /// FIFO empty.
    Empty = 0,
    /// Less than 1/4 full.
    BelowQuarter = 1,
    /// Less than 3/4 full.
    BelowThreeQuarters = 2,
    /// Full but for one sample.
    AlmostFull = 3,
}

/// RX FIFO level at which RXR is set (and the RX interrupt fires).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum RxThreshold {
    /// At least one sample.
    One = 0,
    /// At least 1/4 full.
    Quarter = 1,
    /// At least 3/4 full.
    ThreeQuarters = 2,
    /// Full.
    Full = 3,
}

/// Status flags.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Status(pub u32);

impl Status {
    /// TX FIFO underrun (latched).
    pub fn tx_error(self) -> bool {
        self.0 & CS_TXERR != 0
    }
    /// RX FIFO overrun (latched).
    pub fn rx_error(self) -> bool {
        self.0 & CS_RXERR != 0
    }
    /// TX FIFO holds a whole number of frames.
    pub fn tx_in_sync(self) -> bool {
        self.0 & CS_TXSYNC != 0
    }
    /// RX FIFO holds a whole number of frames.
    pub fn rx_in_sync(self) -> bool {
        self.0 & CS_RXSYNC != 0
    }
    /// TX FIFO empty.
    pub fn tx_empty(self) -> bool {
        self.0 & CS_TXE != 0
    }
}

/// Interrupt sources (INTEN / INTSTC bits).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Interrupts(pub u32);

impl Interrupts {
    /// TX FIFO needs writing (TXW).
    pub const TX: Self = Self(1 << 0);
    /// RX FIFO needs reading (RXR).
    pub const RX: Self = Self(1 << 1);
    /// TX underrun.
    pub const TX_ERROR: Self = Self(1 << 2);
    /// RX overrun.
    pub const RX_ERROR: Self = Self(1 << 3);
}

/// The configured PCM interface.
#[derive(Debug)]
pub struct Pcm<P: ValidPinout> {
    _pcm: PCM,
    pins: P,
    regs: Mmio,
    config: PcmConfig,
}

impl<P: ValidPinout> Pcm<P> {
    /// Configures the interface (stopped) and clears the FIFOs. As master,
    /// the PCM clock must already run, or the FIFO clear cannot complete
    /// and `Err(NoClock)` is returned.
    pub fn new(pcm: PCM, pins: P, config: PcmConfig) -> Result<Self, Error> {
        let mut this = Self {
            _pcm: pcm,
            pins,
            regs: PCM::regs(),
            config,
        };
        this.configure(config)?;
        Ok(this)
    }

    /// Stops the interface and applies `config`.
    pub fn configure(&mut self, config: PcmConfig) -> Result<(), Error> {
        config.validate()?;
        let r = self.regs;
        r.write(CS, 0);
        r.write(MODE, config.mode_bits() | MODE_CLK_DIS);
        r.write(TXC, PcmConfig::channel_bits(&config.tx));
        r.write(RXC, PcmConfig::channel_bits(&config.rx));
        r.write(MODE, config.mode_bits());
        r.write(INTEN, 0);
        r.write(INTSTC, 0xF);
        let sex = if config.rx_sign_extend { CS_RXSEX } else { 0 };
        r.write(CS, CS_EN | CS_STBY | sex);
        self.config = config;
        self.clear_fifos()
    }

    /// Current configuration.
    pub fn config(&self) -> PcmConfig {
        self.config
    }

    /// Stops the interface and returns the pins.
    pub fn free(self) -> (PCM, P) {
        self.regs.write(CS, 0);
        (self._pcm, self.pins)
    }

    fn modify_cs(&mut self, mask: u32, value: u32) {
        // Never write back the W1C error flags or W1SC clears by accident.
        let keep = !(CS_TXERR | CS_RXERR | CS_TXCLR | CS_RXCLR);
        let old = self.regs.read(CS) & keep;
        self.regs.write(CS, (old & !mask) | (value & mask));
    }

    /// Waits two PCM clocks using the SYNC bit.
    pub fn wait_two_clocks(&mut self) -> Result<(), Error> {
        let want = self.regs.read(CS) & CS_SYNC ^ CS_SYNC;
        self.modify_cs(CS_SYNC, want);
        for _ in 0..SYNC_POLLS {
            if self.regs.read(CS) & CS_SYNC == want {
                return Ok(());
            }
        }
        Err(Error::NoClock)
    }

    /// Clears both FIFOs (takes two PCM clocks).
    pub fn clear_fifos(&mut self) -> Result<(), Error> {
        let old = self.regs.read(CS) & !(CS_TXERR | CS_RXERR);
        self.regs.write(CS, old | CS_TXCLR | CS_RXCLR);
        self.wait_two_clocks()
    }

    /// Sets the FIFO thresholds for TXW/RXR.
    pub fn set_thresholds(&mut self, tx: TxThreshold, rx: RxThreshold) {
        self.modify_cs(
            0b11 << CS_TXTHR_SHIFT | 0b11 << CS_RXTHR_SHIFT,
            (tx as u32) << CS_TXTHR_SHIFT | (rx as u32) << CS_RXTHR_SHIFT,
        );
    }

    /// Starts transmitting. Write samples into the FIFO first, or it
    /// underruns right away.
    pub fn start_tx(&mut self) {
        self.modify_cs(CS_TXON, CS_TXON);
    }

    /// Stops transmitting.
    pub fn stop_tx(&mut self) {
        self.modify_cs(CS_TXON, 0);
    }

    /// Starts receiving.
    pub fn start_rx(&mut self) {
        self.modify_cs(CS_RXON, CS_RXON);
    }

    /// Stops receiving.
    pub fn stop_rx(&mut self) {
        self.modify_cs(CS_RXON, 0);
    }

    /// Queues one sample (one channel, or both when packed).
    pub fn write(&mut self, sample: u32) -> nb::Result<(), core::convert::Infallible> {
        if self.regs.read(CS) & CS_TXD == 0 {
            return Err(nb::Error::WouldBlock);
        }
        self.regs.write(FIFO, sample);
        Ok(())
    }

    /// Queues all `samples`, waiting for room.
    pub fn write_blocking(&mut self, samples: &[u32]) {
        for &s in samples {
            nb::block!(self.write(s)).ok();
        }
    }

    /// Reads one sample if available.
    pub fn read(&mut self) -> nb::Result<u32, core::convert::Infallible> {
        if self.regs.read(CS) & CS_RXD == 0 {
            return Err(nb::Error::WouldBlock);
        }
        Ok(self.regs.read(FIFO))
    }

    /// Fills `samples`, waiting for each.
    pub fn read_blocking(&mut self, samples: &mut [u32]) {
        for s in samples {
            *s = nb::block!(self.read()).unwrap_or(0);
        }
    }

    /// Status flags.
    pub fn status(&self) -> Status {
        Status(self.regs.read(CS))
    }

    /// Clears the latched TX/RX FIFO errors.
    pub fn clear_errors(&mut self) {
        let old = self.regs.read(CS) & !(CS_TXCLR | CS_RXCLR);
        self.regs.write(CS, old | CS_TXERR | CS_RXERR);
    }

    /// Enables DMA requests. TX DREQ while fewer than `tx_req` words are
    /// queued, RX DREQ when more than `rx_req` are; the panic levels raise
    /// the AXI priority (reset values: 0x30, 0x20, 0x10, 0x30).
    pub fn enable_dma(&mut self, tx_req: u8, rx_req: u8, tx_panic: u8, rx_panic: u8) {
        self.regs.write(
            DREQ,
            (tx_panic as u32 & 0x7F) << 24
                | (rx_panic as u32 & 0x7F) << 16
                | (tx_req as u32 & 0x7F) << 8
                | rx_req as u32 & 0x7F,
        );
        self.modify_cs(CS_DMAEN, CS_DMAEN);
    }

    /// Disables DMA requests.
    pub fn disable_dma(&mut self) {
        self.modify_cs(CS_DMAEN, 0);
    }

    /// Bus address of the FIFO register, for DMA ([`DREQ_TX`],
    /// [`DREQ_RX`]).
    pub fn fifo_bus_address(&self) -> u32 {
        pac::bus_address(PCM::BASE + FIFO).unwrap()
    }

    /// Enables interrupt sources (VC IRQ 55, `interrupt::Interrupt::Pcm`).
    pub fn enable_interrupts(&mut self, irqs: Interrupts) {
        self.regs.set_bits(INTEN, irqs.0);
    }

    /// Disables interrupt sources.
    pub fn disable_interrupts(&mut self, irqs: Interrupts) {
        self.regs.clear_bits(INTEN, irqs.0);
    }

    /// Pending interrupt sources.
    pub fn pending_interrupts(&self) -> Interrupts {
        Interrupts(self.regs.read(INTSTC))
    }

    /// Clears pending interrupt sources.
    pub fn clear_interrupts(&mut self, irqs: Interrupts) {
        self.regs.write(INTSTC, irqs.0);
    }

    /// PDM input mode (MODE.PDME): channel 1 of the receiver takes a PDM
    /// microphone stream on PCM_DIN and decimates it by 16, or by 32 with
    /// `decimate_by_32` (MODE.PDMN); bits per Broadcom's `pcm.h`
    /// (`PCM_MODE_A_PDME`/`PDMN`), behaviour per the BCM2711 datasheet
    /// 7.7. Call while stopped.
    pub fn set_pdm_input(&mut self, enable: bool, decimate_by_32: bool) {
        let bits = if enable { MODE_PDME } else { 0 } | if decimate_by_32 { MODE_PDMN } else { 0 };
        self.regs.modify(MODE, MODE_PDME | MODE_PDMN, bits);
    }

    /// Gray code input mode (BCM2711 datasheet 7.8, `PCM_GRAY`): the
    /// receiver decodes a gray-coded input instead of PCM frames. Enabling
    /// also clears the gray logic.
    pub fn set_gray_mode(&mut self, enable: bool) {
        self.regs
            .write(GRAY, if enable { GRAY_EN | GRAY_CLR } else { GRAY_CLR });
    }

    /// Pushes the partly filled gray-mode RX buffer into the RX FIFO.
    pub fn gray_flush(&mut self) {
        self.regs.set_bits(GRAY, GRAY_FLUSH);
    }

    /// Gray mode state: (RX FIFO level, bits flushed last time, RX buffer
    /// fill level), from `PCM_GRAY` bits 21:16, 15:10, 9:4.
    pub fn gray_status(&self) -> (u8, u8, u8) {
        let g = self.regs.read(GRAY);
        (
            ((g >> 16) & 0x3F) as u8,
            ((g >> 10) & 0x3F) as u8,
            ((g >> 4) & 0x3F) as u8,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn channel_bits() {
        // 16-bit at position 1: WID = 8, POS = 1, EN.
        let c = ChannelConfig {
            position: 1,
            width: 16,
        };
        assert_eq!(c.bits(), 1 << 14 | 1 << 4 | 8);
        // 32-bit needs the width extension: 32 - 8 = 24 = 16 + 8.
        let c = ChannelConfig {
            position: 33,
            width: 32,
        };
        assert_eq!(c.bits(), 1 << 15 | 1 << 14 | 33 << 4 | 8);
        let c = ChannelConfig {
            position: 0,
            width: 8,
        };
        assert_eq!(c.bits(), 1 << 14);
    }

    #[test]
    fn i2s_mode() {
        let cfg = PcmConfig::i2s(16, 32);
        // FLEN = 63, FSLEN = 32, CLKI, FSI, masters.
        assert_eq!(cfg.mode_bits(), 63 << 10 | 32 | MODE_CLKI | MODE_FSI);
        assert_eq!(cfg.validate(), Ok(()));
        let txc = PcmConfig::channel_bits(&cfg.tx);
        assert_eq!(txc >> 16, (1 << 14 | 1 << 4 | 8));
        assert_eq!(txc & 0xFFFF, (1 << 14 | 33 << 4 | 8));
        assert_eq!(
            PcmConfig::i2s_slave(16, 32).mode_bits() & (MODE_CLKM | MODE_FSM),
            MODE_CLKM | MODE_FSM
        );
    }

    #[test]
    fn validation() {
        let mut cfg = PcmConfig::i2s(16, 32);
        cfg.tx[0] = Some(ChannelConfig {
            position: 0,
            width: 33,
        });
        assert_eq!(cfg.validate(), Err(Error::BadChannel));
        cfg = PcmConfig::i2s(16, 32);
        cfg.frame_length = 0;
        assert_eq!(cfg.validate(), Err(Error::BadFrame));
    }
}

//! RNG200 hardware random number generator.
//!
//! The BCM2711 RNG is Broadcom's iProc RNG200 (`brcm,bcm2711-rng200`); it is
//! not in the BCM2711 datasheet. Register layout, start-up and error
//! recovery follow Linux' `iproc-rng200.c` and the Raspberry Pi kernel's
//! BCM2711 additions (bit-count threshold, sample rate, warm-up).
//!
//! The generator is a true random number generator with health tests (a
//! NIST failure or a lock-up triggers a reset here). Linux feeds it into the
//! kernel entropy pool rather than using it directly; [`Rng`] implements
//! [`rand_core::CryptoRng`] on that basis, but for keys prefer seeding a
//! CSPRNG (e.g. ChaCha) from it over using it raw.
//!
//! ```no_run
//! # use bcm2711_hal::{pac::Peripherals, rng::Rng};
//! let p = Peripherals::take().unwrap();
//! let mut rng = Rng::new(p.RNG);
//! let x = rng.next_u32().unwrap();
//! ```

use crate::arch_timer;
use crate::pac::{Mmio, Peripheral, RNG};

const RNG_CTRL: usize = 0x00;
const RNG_SOFT_RESET: usize = 0x04;
const RBG_SOFT_RESET: usize = 0x08;
const TOTAL_BIT_COUNT: usize = 0x0C;
const TOTAL_BIT_COUNT_THRESHOLD: usize = 0x10;
const INT_STATUS: usize = 0x18;
const FIFO_DATA: usize = 0x20;
const FIFO_COUNT: usize = 0x24;

const CTRL_RBGEN_MASK: u32 = 0x1FFF;
const CTRL_RBGEN_ENABLE: u32 = 0x1;
/// Sample rate field (Raspberry Pi kernel: 3 = 1 MHz).
const CTRL_SAMPLE_RATE: u32 = 0x3 << 13;
const SOFT_RESET: u32 = 0x1;
const INT_MASTER_FAIL_LOCKUP: u32 = 0x8000_0000;
const INT_NIST_FAIL: u32 = 0x20;
const FIFO_COUNT_MASK: u32 = 0xFF;
/// FIFO threshold field of FIFO_COUNT (bits 15:8).
const FIFO_THRESHOLD_SHIFT: u32 = 8;
/// Bits discarded after start-up (the first numbers are less random).
const WARMUP_BITS: u32 = 0x40000;

/// How long to wait for data before giving up.
const TIMEOUT_MS: u64 = 100;

/// Errors of the RNG.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// No data within 100 ms (generator not running).
    Timeout,
}

/// The hardware RNG.
#[derive(Debug)]
pub struct Rng {
    _rng: RNG,
    regs: Mmio,
    /// Number of resets after health-test failures.
    resets: u32,
}

impl Rng {
    /// Takes and starts the RNG. The first numbers become available after
    /// the warm-up (a fraction of a second).
    pub fn new(rng: RNG) -> Self {
        let mut this = Self {
            _rng: rng,
            regs: RNG::regs(),
            resets: 0,
        };
        this.start();
        this
    }

    fn start(&mut self) {
        let r = self.regs;
        if r.read(RNG_CTRL) & CTRL_RBGEN_MASK != 0 {
            // Already running (e.g. started by the firmware or a previous
            // program): keep it.
            return;
        }
        r.write(TOTAL_BIT_COUNT_THRESHOLD, WARMUP_BITS);
        r.write(FIFO_COUNT, 2 << FIFO_THRESHOLD_SHIFT);
        // As bcm2711_rng200_init: the whole RBGEN field, not just bit 0.
        r.write(RNG_CTRL, CTRL_SAMPLE_RATE | CTRL_RBGEN_MASK);
    }

    /// Resets the generator after a health-test failure, as Linux'
    /// `iproc_rng200_restart`.
    fn restart(&mut self) {
        let r = self.regs;
        r.write(RNG_CTRL, r.read(RNG_CTRL) & !CTRL_RBGEN_MASK);
        r.write(INT_STATUS, 0xFFFF_FFFF);
        r.write(RBG_SOFT_RESET, r.read(RBG_SOFT_RESET) | SOFT_RESET);
        r.write(RNG_SOFT_RESET, r.read(RNG_SOFT_RESET) | SOFT_RESET);
        r.write(RNG_SOFT_RESET, r.read(RNG_SOFT_RESET) & !SOFT_RESET);
        r.write(RBG_SOFT_RESET, r.read(RBG_SOFT_RESET) & !SOFT_RESET);
        r.write(
            RNG_CTRL,
            (r.read(RNG_CTRL) & !CTRL_RBGEN_MASK) | CTRL_RBGEN_ENABLE,
        );
        self.resets += 1;
    }

    /// Number of resets after health-test failures since [`Rng::new`].
    pub fn resets(&self) -> u32 {
        self.resets
    }

    /// Words waiting in the FIFO.
    pub fn available(&self) -> u32 {
        self.regs.read(FIFO_COUNT) & FIFO_COUNT_MASK
    }

    /// Whether the warm-up is over.
    pub fn is_ready(&self) -> bool {
        self.regs.read(TOTAL_BIT_COUNT) > 16
    }

    /// One random word if one is ready.
    pub fn try_next_u32(&mut self) -> Option<u32> {
        let r = self.regs;
        if r.read(INT_STATUS) & (INT_MASTER_FAIL_LOCKUP | INT_NIST_FAIL) != 0 {
            self.restart();
            return None;
        }
        if !self.is_ready() || self.available() == 0 {
            return None;
        }
        Some(r.read(FIFO_DATA))
    }

    /// One random word, waiting up to 100 ms.
    pub fn next_u32(&mut self) -> Result<u32, Error> {
        let start = arch_timer::now();
        loop {
            if let Some(v) = self.try_next_u32() {
                return Ok(v);
            }
            if arch_timer::now() - start > arch_timer::Duration::millis(TIMEOUT_MS) {
                return Err(Error::Timeout);
            }
            core::hint::spin_loop();
        }
    }

    /// Fills `dest` with random bytes.
    pub fn fill(&mut self, dest: &mut [u8]) -> Result<(), Error> {
        for chunk in dest.chunks_mut(4) {
            let w = self.next_u32()?.to_le_bytes();
            chunk.copy_from_slice(&w[..chunk.len()]);
        }
        Ok(())
    }
}

impl rand_core::RngCore for Rng {
    /// Panics if the generator does not deliver within 100 ms; use
    /// [`Rng::next_u32`] or `try_fill_bytes` to handle that.
    fn next_u32(&mut self) -> u32 {
        Rng::next_u32(self).expect("RNG200 timeout")
    }

    fn next_u64(&mut self) -> u64 {
        let lo = rand_core::RngCore::next_u32(self) as u64;
        let hi = rand_core::RngCore::next_u32(self) as u64;
        hi << 32 | lo
    }

    fn fill_bytes(&mut self, dest: &mut [u8]) {
        self.fill(dest).expect("RNG200 timeout")
    }

    fn try_fill_bytes(&mut self, dest: &mut [u8]) -> Result<(), rand_core::Error> {
        self.fill(dest).map_err(|_| {
            rand_core::Error::from(
                core::num::NonZeroU32::new(rand_core::Error::CUSTOM_START).unwrap(),
            )
        })
    }
}

impl rand_core::CryptoRng for Rng {}

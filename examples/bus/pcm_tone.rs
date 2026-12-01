//! Plays a 1 kHz sine tone over I2S: 48 kHz, 16-bit stereo in 32-bit slots,
//! master, on GPIO18 (BCLK), 19 (LRCLK) and 21 (DOUT). Connect an I2S DAC
//! such as a PCM5102A. The bit clock (3.072 MHz) comes from PLLD_PER via
//! the PCM clock generator with a 1-stage MASH.

#![no_std]
#![no_main]

use bcm2711_hal::clocks::{ClockId, ClockManager, ClockSource, Mash};
use bcm2711_hal::fugit::RateExtU32;
use bcm2711_hal::pcm::{NoPin, Pcm, PcmConfig};
use bcm2711_hal::{self as hal, entry, pac};
use panic_halt as _;

entry!(main);

/// One period of a 1 kHz sine at 48 kHz (48 samples), amplitude 1/4 full
/// scale, precomputed so no floating-point math is needed.
const SINE: [i16; 48] = [
    0, 1069, 2120, 3135, 4096, 4987, 5793, 6500, 7094, 7568, 7913, 8122, 8192, 8122, 7913, 7568,
    7094, 6500, 5793, 4987, 4096, 3135, 2120, 1069, 0, -1069, -2120, -3135, -4096, -4987, -5793,
    -6500, -7094, -7568, -7913, -8122, -8192, -8122, -7913, -7568, -7094, -6500, -5793, -4987,
    -4096, -3135, -2120, -1069,
];

fn main() -> ! {
    let p = pac::Peripherals::take().unwrap();
    let pins = hal::gpio::Pins::new(p.GPIO);

    // 48 kHz * 2 slots * 32 bits = 3.072 MHz.
    let mut cm = ClockManager::new(p.CM);
    cm.enable(
        ClockId::Pcm,
        ClockSource::PlldPer,
        3_072.kHz(),
        Mash::Stage1,
    )
    .unwrap();

    let pins = (
        pins.gpio18.into_alt0(),
        pins.gpio19.into_alt0(),
        NoPin,
        pins.gpio21.into_alt0(),
    );
    let mut pcm = Pcm::new(p.PCM, pins, PcmConfig::i2s(16, 32)).unwrap();

    // Preload a frame, then keep the FIFO fed.
    pcm.write_blocking(&[0, 0]);
    pcm.start_tx();
    loop {
        for &s in SINE.iter() {
            let s = s as i32 as u32;
            pcm.write_blocking(&[s, s]);
        }
        if pcm.status().tx_error() {
            pcm.clear_errors();
        }
    }
}
